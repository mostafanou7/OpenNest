# AWS Deployment

This deploys OpenNest Web as one Linux container on ECS Fargate:

- ASP.NET Core UI/API
- `nest_physics.so`
- `nfp_nest.so`
- public Application Load Balancer

## Prerequisites

- AWS CLI authenticated to the target account
- Docker Desktop or Docker Engine
- Permissions for ECR, ECS, EC2/VPC, IAM, CloudFormation, CloudWatch Logs, and ELB

## One-command Deploy

From the repository root:

```powershell
.\deploy\aws\deploy.ps1 -Region us-east-1 -StackName opennest-web
```

The script will:

1. Create an ECR repository if needed.
2. Build the Linux `amd64` Docker image.
3. Push the image to ECR.
4. Deploy or update the ECS Fargate stack.
5. Print the public load balancer URL.

## Cost Note

The stack creates always-on AWS resources: Fargate task, Application Load Balancer, VPC networking, and logs.
Delete the stack when not testing:

```powershell
aws cloudformation delete-stack --stack-name opennest-web --region us-east-1
```

ECR images are not deleted by the CloudFormation stack. Remove them separately if desired.
