param(
    [string]$Region = "us-east-1",
    [string]$StackName = "opennest-web",
    [string]$RepositoryName = "opennest-web",
    [string]$ImageTag = "latest",
    [string]$ServiceName = "opennest-web",
    [string]$Cpu = "1024",
    [string]$Memory = "2048",
    [int]$DesiredCount = 1
)

$ErrorActionPreference = "Stop"

function Require-Command($Name) {
    if (-not (Get-Command $Name -ErrorAction SilentlyContinue)) {
        throw "Required command '$Name' was not found on PATH."
    }
}

Require-Command aws
Require-Command docker

$repoRoot = Resolve-Path (Join-Path $PSScriptRoot "..\..")
$accountId = aws sts get-caller-identity --query Account --output text
$registry = "$accountId.dkr.ecr.$Region.amazonaws.com"
$repositoryUri = "$registry/$RepositoryName"
$imageUri = "$repositoryUri`:$ImageTag"

Write-Host "Ensuring ECR repository $RepositoryName exists in $Region..."
aws ecr describe-repositories --repository-names $RepositoryName --region $Region *> $null
if ($LASTEXITCODE -ne 0) {
    aws ecr create-repository --repository-name $RepositoryName --region $Region | Out-Null
}

Write-Host "Logging Docker into ECR..."
aws ecr get-login-password --region $Region | docker login --username AWS --password-stdin $registry

Write-Host "Building Linux container image $imageUri..."
docker build --platform linux/amd64 -t $imageUri $repoRoot

Write-Host "Pushing $imageUri..."
docker push $imageUri

Write-Host "Deploying CloudFormation stack $StackName..."
aws cloudformation deploy `
    --region $Region `
    --stack-name $StackName `
    --template-file (Join-Path $PSScriptRoot "ecs-fargate.yml") `
    --capabilities CAPABILITY_IAM `
    --parameter-overrides `
        ServiceName=$ServiceName `
        ContainerImage=$imageUri `
        Cpu=$Cpu `
        Memory=$Memory `
        DesiredCount=$DesiredCount

Write-Host "Deployment outputs:"
aws cloudformation describe-stacks `
    --region $Region `
    --stack-name $StackName `
    --query "Stacks[0].Outputs" `
    --output table
